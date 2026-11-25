cmake_minimum_required(VERSION 3.16)
project(ignition_sensors_vendor VERSION 6.9.0)

find_package(ament_cmake REQUIRED)
# This single-component overlay uses the installed Fortress base ABI. A base
# upgrade needs an explicit source update and native qualification, not a
# silently rebuilt 6.9.0 implementation against different private layouts.
find_package(ignition-sensors6 6.9.0 EXACT REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(SENSOR REQUIRED ignition-sensors6-gpu_lidar)
list(REMOVE_ITEM SENSOR_LIBRARIES ignition-sensors6-gpu_lidar)

add_library(ignition-sensors6-gpu_lidar SHARED GpuLidarSensor.cc)
target_compile_features(ignition-sensors6-gpu_lidar PRIVATE cxx_std_17)
target_include_directories(ignition-sensors6-gpu_lidar PRIVATE ${SENSOR_INCLUDE_DIRS})
target_compile_options(ignition-sensors6-gpu_lidar PRIVATE ${SENSOR_CFLAGS_OTHER})
target_link_directories(ignition-sensors6-gpu_lidar PRIVATE ${SENSOR_LIBRARY_DIRS})
target_link_libraries(ignition-sensors6-gpu_lidar PRIVATE ${SENSOR_LIBRARIES}
  ignition-sensors6-lidar ignition-sensors6-rendering ignition-common4-events)
target_link_options(ignition-sensors6-gpu_lidar PRIVATE -Wl,-z,defs)
set_target_properties(ignition-sensors6-gpu_lidar PROPERTIES
  VERSION 6.9.0 SOVERSION 6)
install(TARGETS ignition-sensors6-gpu_lidar LIBRARY DESTINATION lib)
install(FILES PROVENANCE.md LICENSE upstream_files.json indexed-angles.patch
  DESTINATION share/${PROJECT_NAME})
ament_environment_hooks("env/sensor.dsv.in")
ament_package()
