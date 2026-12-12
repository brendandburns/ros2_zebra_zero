cmake_minimum_required(VERSION 3.10)
project(zebra_zero)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

find_path(NMC_INCLUDE_DIR NAMES nmc/driver.h)
find_library(NMC_LIBRARY NAMES newnmc)
if(NOT NMC_INCLUDE_DIR OR NOT EXISTS "${NMC_INCLUDE_DIR}/nmc/driver.h"
   OR NOT NMC_LIBRARY OR NOT EXISTS "${NMC_LIBRARY}")
  message(FATAL_ERROR
    "NMC not found. Install its headers and libnewnmc, or set NMC_INCLUDE_DIR and NMC_LIBRARY.")
endif()

set(DEPS
  pluginlib
  rcpputils
  hardware_interface
  controller_interface
  realtime_tools
  trajectory_msgs
  rclcpp
)

# Uncomment this to run with a mock robot.
# add_definitions(-DMOCK_HARDWARE)

foreach(Dependency IN ITEMS ${DEPS})
  find_package(${Dependency} REQUIRED)
endforeach()

add_library(
    zebra_zero
    SHARED
    src/mock.cpp
    src/nmc.cpp
    src/servo.cpp
    src/hal.cpp
    src/mock-hal.cpp
    src/real-hal.cpp
    src/hardware.cpp
    src/controller.cpp
)
target_include_directories(zebra_zero
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include/zebra_zero>
  PRIVATE
    ${NMC_INCLUDE_DIR}
)
#ament_target_dependencies(zebra_zero PUBLIC ${DEPS})
target_link_libraries(zebra_zero
  PRIVATE ${NMC_LIBRARY}
  PUBLIC rclcpp::rclcpp hardware_interface::hardware_interface controller_interface::controller_interface
)

find_package(rclcpp REQUIRED)
add_executable(zebra_zero_node
               src/zebra_zero_node.cpp)
target_link_libraries(zebra_zero_node PRIVATE rclcpp::rclcpp)
#ament_target_dependencies(zebra_zero_node rclcpp)

pluginlib_export_plugin_description_file(hardware_interface zebra_zero.xml)
pluginlib_export_plugin_description_file(controller_interface zebra_zero.xml)

install(TARGETS
  zebra_zero_node 
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch config urdf
  DESTINATION share/zebra_zero
)

install(
  DIRECTORY include/
  DESTINATION include/zebra_zero
)

# install(
#  DIRECTORY description/launch description/ros2_control description/urdf
#  DESTINATION share/ros2_control_demo_example_7
#)

# install(
#     TARGETS send_trajectory
#     RUNTIME DESTINATION lib/ros2_control_demo_example_7
#)

install(TARGETS zebra_zero
  EXPORT zebra_zero
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_hardware test/test_hardware.cpp)
  target_link_libraries(test_hardware zebra_zero)

  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_targets(zebra_zero HAS_LIBRARY_TARGET)
ament_export_dependencies(${DEPS})
ament_package()
