cmake_minimum_required(VERSION 3.8)
project(luggage_gazebo)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

find_package(ignition-gazebo6 REQUIRED)
add_executable(rigid_attachment_probe src/rigid_attachment_probe.cpp)
target_compile_features(rigid_attachment_probe PRIVATE cxx_std_17)
target_link_libraries(rigid_attachment_probe ignition-gazebo6::ignition-gazebo6)
install(TARGETS rigid_attachment_probe DESTINATION lib/${PROJECT_NAME})

ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY launch worlds models config rviz
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/pickup_box_spawner_node.py
  scripts/depth_image_republisher.py
  scripts/camera_info_alias.py
  scripts/mid360_scan_pattern_node.py
  scripts/scene_viz_node.py
  scripts/pick_retreat_eval_driver.py
  scripts/place_smoke_driver.py
  scripts/pack_eval_driver.py
  scripts/place_only_eval_driver.py
  scripts/cargo_map_integrate_eval_driver.py
  scripts/motion_occ_eval_driver.py
  scripts/m3_three_box_driver.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(native_attachment_controls_pytest test/test_native_attachment_controls.py)
  ament_add_pytest_test(rigid_attachment_pytest test/test_rigid_attachment.py)
  ament_add_pytest_test(attachment_worker_pytest test/test_attachment_worker.py)
  ament_add_pytest_test(pose_text_pytest test/test_pose_text.py)
  ament_add_pytest_test(frame_migration_tools_pytest test/test_frame_migration_tools.py)
  ament_add_pytest_test(rehearsal_evidence_pytest test/test_rehearsal_evidence.py)
  ament_add_pytest_test(eval_metrics_pytest test/test_eval_metrics.py)
  ament_add_pytest_test(wait_yolo_boxes_ring_pytest test/test_wait_yolo_boxes_ring.py)
  ament_add_pytest_test(yolo_not_ready_dump_identity_pytest test/test_yolo_not_ready_dump_identity.py)
  ament_add_pytest_test(place_metrics_pytest test/test_place_metrics.py)
  ament_add_pytest_test(place_gt_dump_pytest test/test_place_gt_dump.py)
  ament_add_pytest_test(sim_livox_bridge_pytest test/test_sim_livox_bridge.py)
  ament_add_pytest_test(mid360_scan_pattern_pytest test/test_mid360_scan_pattern.py)
  ament_add_pytest_test(depth_image_republisher_pytest test/test_depth_image_republisher.py)
  ament_add_pytest_test(dsim2_observe_geometry_pytest test/test_dsim2_observe_geometry.py)
  ament_add_pytest_test(place_only_fixture_pytest test/test_place_only_fixture.py)
  ament_add_pytest_test(carry_transition_pytest test/test_carry_transition.py)
  ament_add_pytest_test(m3_place_event_order_pytest test/test_m3_place_event_order.py)
  ament_add_pytest_test(simulation_release_pytest test/test_simulation_release.py)
  # launch_testing otherwise imports unrelated sibling suites during discovery.
  foreach(suite operation_entry_survey operation_initialization)
    ament_add_pytest_test(${suite}_pytest test/test_${suite}.py
      ENV "PYTEST_DISABLE_PLUGIN_AUTOLOAD=1"
      APPEND_ENV "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/../luggage_planning/test")
  endforeach()
  foreach(suite lidar_evidence uld_scan_audit)
    ament_add_pytest_test(${suite}_pytest "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/production/test_${suite}.py"
      ENV "PYTEST_DISABLE_PLUGIN_AUTOLOAD=1" TIMEOUT 180)
  endforeach()
endif()

# Export the GZ_SIM_RESOURCE_PATH entry so model:// URIs in the world and
# package:// URIs inside the robot URDF resolve inside Gazebo Fortress.
ament_environment_hooks("env/${PROJECT_NAME}.dsv.in")

ament_package()
