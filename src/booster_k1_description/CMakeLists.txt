cmake_minimum_required(VERSION 3.20)
project(booster_k1_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config meshes mjcf urdf
  DESTINATION share/${PROJECT_NAME}
)

install(
  FILES LICENSE_booster_assets
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
