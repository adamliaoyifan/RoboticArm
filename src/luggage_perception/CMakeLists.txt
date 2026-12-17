cmake_minimum_required(VERSION 3.8)
project(luggage_perception)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# The O ray adapters share one acquisition-time, actual-URDF self mask.
find_package(rclcpp REQUIRED)
find_package(luggage_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_perception REQUIRED)
find_package(GLUT REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(urdf REQUIRED)
find_package(srdfdom REQUIRED)
find_package(OpenSSL REQUIRED)
find_package(yaml-cpp REQUIRED)
add_library(lidar_frontend STATIC src/lidar_admission_and_filter.cpp src/lidar_fk_deskew.cpp src/lidar_noise_filter.cpp src/lidar_imu_tier1.cpp)
target_compile_features(lidar_frontend PUBLIC cxx_std_17)
target_include_directories(lidar_frontend PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
ament_target_dependencies(lidar_frontend moveit_core)
target_link_libraries(lidar_frontend yaml-cpp)
add_executable(observer_self_mask_node src/observer_self_mask_node.cpp)
# Link ShapeMask only. The package export also pulls moveit_semantic_world,
# whose interface lists OpenCV contrib modules this Jetson's OpenCV 4.8
# dev package does not ship. The node includes shape_mask.h and nothing else
# from moveit_ros_perception.
ament_target_dependencies(observer_self_mask_node rclcpp moveit_core
  sensor_msgs std_msgs tf2_ros urdf srdfdom luggage_msgs)
target_link_libraries(observer_self_mask_node
  moveit_ros_perception::moveit_point_containment_filter
  OpenSSL::Crypto lidar_frontend)
target_compile_options(observer_self_mask_node PRIVATE -Wall -Wextra)
install(TARGETS observer_self_mask_node DESTINATION lib/${PROJECT_NAME})

# NOTE: ament_python_install_package COPIES the package under
# install/*/dist-packages (the scripts below stay symlinks only under
# --symlink-install). Library edits are invisible to installed CLIs until
# `colcon build --packages-select luggage_perception` reruns; the eval
# CLIs guard this with --check-install (eval/run_provenance.py).
ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

# Canonical external assets; override for standalone package builds.
set(LUGGAGE_SEMANTIC_VENDOR_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../third_party/perception/vendor"
  CACHE PATH "Offline YOLO/CLIP source assets")
# YOLO-World checkpoint. Optional until scripts/download_yolo_world.sh runs.
if(EXISTS "${LUGGAGE_SEMANTIC_VENDOR_DIR}/yolov8s-world.pt")
  install(FILES "${LUGGAGE_SEMANTIC_VENDOR_DIR}/yolov8s-world.pt"
    DESTINATION share/${PROJECT_NAME}/models)
else()
  message(WARNING "yolov8s-world.pt missing; run scripts/download_yolo_world.sh before semantic bringup")
endif()

# Offline CLIP vendor (package + deps + ViT-B/32 weights) so YOLO-World
# backends never trigger ultralytics' network auto-install. Search order in
# semantic_segmenter._setup_clip_vendor: $LUGGAGE_CLIP_VENDOR_DIR, source
# tree, this share location.
install(DIRECTORY "${LUGGAGE_SEMANTIC_VENDOR_DIR}/"
  DESTINATION share/${PROJECT_NAME}/vendor
  PATTERN "yolov8s-world.pt" EXCLUDE
  PATTERN ".git" EXCLUDE
  PATTERN "__pycache__" EXCLUDE
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(xacro REQUIRED)
  execute_process(COMMAND /usr/bin/python3
    ${CMAKE_CURRENT_SOURCE_DIR}/test/generate_lidar_test_robot.py
    ${CMAKE_CURRENT_SOURCE_DIR}/.. ${CMAKE_CURRENT_BINARY_DIR}/lidar_test_robot.urdf
    COMMAND_ERROR_IS_FATAL ANY)
  ament_add_gtest(test_lidar_frontend test/test_lidar_frontend.cpp)
  target_link_libraries(test_lidar_frontend lidar_frontend)
  ament_target_dependencies(test_lidar_frontend urdf srdfdom)
  target_compile_definitions(test_lidar_frontend PRIVATE
    LIDAR_TEST_URDF="${CMAKE_CURRENT_BINARY_DIR}/lidar_test_robot.urdf"
    LIDAR_TEST_SRDF="${CMAKE_CURRENT_SOURCE_DIR}/../elfin_moveit_config/config/S20.srdf")
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(luggage_perception_pytest test TIMEOUT 300)
endif()

install(PROGRAMS
  scripts/observer_depth_node.py
  scripts/observer_lidar_node.py
  scripts/calibrate_lidar_structure.py
  scripts/cargo_observation_node.py
  scripts/luggage_detector_node.py
  scripts/sensor_preprocessor_node.py
  scripts/pickup_pipeline_node.py
  scripts/d555_transport_adapter_node.py
  scripts/semantic_segmenter_node.py
  scripts/semantic_point_filter_node.py
  scripts/cargo_volume_mapper_node.py
  scripts/dump_camera_frames.py
  scripts/handeye_capture.py
  scripts/handeye_solve.py
  scripts/pendant_bag_replay_eval.py
  scripts/backfill_pickup_labels.py
  scripts/export_lidar_camera_calib.py
  scripts/table_patch_icp.py
  scripts/viz_eef_tf_fit.py
  scripts/perception_site.sh
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
