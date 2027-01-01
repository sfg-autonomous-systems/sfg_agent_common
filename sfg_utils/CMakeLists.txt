cmake_minimum_required(VERSION 3.20)
project(sfg_utils)

include("cmake/add_library.cmake")
include("cmake/generate_python_stubs.cmake")

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ########################################################################################################
# Find dependencies.                                                                                     #
# ########################################################################################################
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(magic_enum CONFIG REQUIRED)
find_package(Python3 COMPONENTS Interpreter Development REQUIRED)
find_package(pybind11 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rmw REQUIRED)

# ########################################################################################################
# Add nodes and libraries.                                                                               #
# ########################################################################################################
set(target_name_cpp "${PROJECT_NAME}")
sfg_utils__add_library("${target_name_cpp}"
  SOURCES
  "src/fqn/ros_fqn_builder.cpp"
  "src/agent_utils.cpp"
  "src/ros_utils.cpp"
  "src/cpp_utils.cpp"
  DEPENDENCIES
  PUBLIC
  rclcpp::rclcpp
  magic_enum::magic_enum
  PRIVATE
  rmw::rmw
)

set(target_name_py "${PROJECT_NAME}_py")
pybind11_add_module("${target_name_py}" MODULE "src/python_bindings.cpp")
target_link_libraries("${target_name_py}" PRIVATE
  "${target_name_cpp}"
)
ament_python_install_package(${PROJECT_NAME})
install(
  TARGETS "${target_name_py}"
  DESTINATION "${PYTHON_INSTALL_DIR}/${PROJECT_NAME}"
)
generate_python_stubs("${target_name_py}"
  OUTPUT_DIRECTORY "${PROJECT_NAME}"
  STUBGEN_ARGS "--enum-class-locations" "RosFqnSegment:${target_name_py}.fqn"
)

install(PROGRAMS
  "sfg_utils/onshape/export.py"
  DESTINATION "lib/${PROJECT_NAME}"
  RENAME "onshape_export"
)

# ########################################################################################################
# Add other files/directories.                                                                           #
# ########################################################################################################
install(DIRECTORY
  "cmake"
  DESTINATION "share/${PROJECT_NAME}/"
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  # The following line skips the linter which checks for copyrights.
  # Comment the line when a copyright and license is added to all source files.
  set(ament_cmake_copyright_FOUND TRUE)

  ament_add_gtest(test_ros_fqn_builder "test/test_ros_fqn_builder.cpp")
  target_link_libraries(test_ros_fqn_builder "${target_name_cpp}")

  ament_add_pytest_test(test_launch_utils "test/test_launch_utils.py")

  # The following line skips cpplint (only works in a git repo).
  # Comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files.
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package(CONFIG_EXTRAS "cmake/common.cmake")