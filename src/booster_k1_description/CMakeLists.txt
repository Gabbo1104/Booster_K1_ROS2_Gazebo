cmake_minimum_required(VERSION 3.20)
project(booster_k1_description)

find_package(ament_cmake REQUIRED)

set(INSTALLED_CONTROLLERS_YAML
  "${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/config/ros2_controllers.yaml"
)
configure_file(
  cm_params_files.yaml.in
  "${CMAKE_CURRENT_BINARY_DIR}/cm_params_files.yaml"
  @ONLY
)

install(
  DIRECTORY config meshes mjcf urdf
  DESTINATION share/${PROJECT_NAME}
)

install(
  FILES
    LICENSE_booster_assets
    "${CMAKE_CURRENT_BINARY_DIR}/cm_params_files.yaml"
  DESTINATION share/${PROJECT_NAME}
)

ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/booster_k1_description.dsv.in")

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
