cmake_minimum_required(VERSION 3.16)
project(ignition_rendering_vendor)

find_package(ament_cmake REQUIRED)
find_program(PATCH_EXECUTABLE patch REQUIRED)
include(ExternalProject)

# Keep the upstream core and its Ogre plugin together. The distro core searches
# its compiled-in plugin directory before IGN_RENDERING_PLUGIN_PATH.
set(rendering_prefix "${CMAKE_INSTALL_PREFIX}/opt/ignition-rendering6")
set(rendering_stage "${CMAKE_CURRENT_BINARY_DIR}/stage")
ExternalProject_Add(rendering
  URL "${CMAKE_CURRENT_SOURCE_DIR}/ignition-rendering6-6.6.4-core-ogre.tar.gz"
  URL_HASH SHA256=a035e3edd49510ae6c444bfdc3d38d8820fa938c2055ffde788eed0c26acb0d8
  UPDATE_COMMAND ""
  PATCH_COMMAND ${PATCH_EXECUTABLE} -p1 --forward -i
    "${CMAKE_CURRENT_SOURCE_DIR}/patches/last-ray.patch"
  COMMAND ${PATCH_EXECUTABLE} -p1 --forward -i
    "${CMAKE_CURRENT_SOURCE_DIR}/patches/startup-canvas.patch"
  COMMAND ${PATCH_EXECUTABLE} -p1 --forward -i
    "${CMAKE_CURRENT_SOURCE_DIR}/patches/planar-rays.patch"
  # Documentation is not shipped in the source subset. Upstream's configure
  # unconditionally copies this directory even when no docs target is built.
  COMMAND ${CMAKE_COMMAND} -E make_directory <SOURCE_DIR>/tutorials/img
  CMAKE_ARGS
    -DCMAKE_INSTALL_PREFIX=${rendering_prefix}
    -DCMAKE_BUILD_TYPE=Release
    -DBUILD_TESTING=OFF
    -DSKIP_ogre2=ON
    -DSKIP_optix=ON
    -DCMAKE_DISABLE_FIND_PACKAGE_IgnOGRE2=ON
  BUILD_COMMAND ${CMAKE_COMMAND} --build <BINARY_DIR>
    --target ignition-rendering6-ogre --parallel 4
  INSTALL_COMMAND ${CMAKE_COMMAND} -E env DESTDIR=${rendering_stage}
    ${CMAKE_COMMAND} --install <BINARY_DIR>
)

# Compile paths for the final prefix, stage the install, then let colcon own
# the final copy. No network fetch, system overwrite or manual link is needed.
install(DIRECTORY "${rendering_stage}${rendering_prefix}/"
  DESTINATION opt/ignition-rendering6 USE_SOURCE_PERMISSIONS)
install(FILES PROVENANCE.md LICENSE upstream_files.json
  DESTINATION share/${PROJECT_NAME})
ament_environment_hooks("env/renderer.dsv.in")
ament_package()
