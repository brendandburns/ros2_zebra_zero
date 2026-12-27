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

include_directories(
  include
)

option(ZEBRA_ZERO_BUILD_REAL_HARDWARE "Build the serial NMC hardware backend" ON)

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

#add_library(nmc
#            SHARED
#            libnmc/nmccom.cpp
#            libnmc/picio.cpp
#            libnmc/picservo.cpp
#            libnmc/picstep.cpp
#            libnmc/sio_util.cpp
#            )
# add_library(nmc STATIC IMPORTED)
# set_target_properties(nmc PROPERTIES IMPORTED_LOCATION /usr/local/lib/libnmc.so)

set(ZEBRA_ZERO_SOURCES
  src/mock.cpp
  src/nmc.cpp
  src/servo.cpp
  src/hal.cpp
  src/mock-hal.cpp
  src/hardware.cpp
  src/controller.cpp
)

add_library(zebra_zero SHARED ${ZEBRA_ZERO_SOURCES})
#ament_target_dependencies(zebra_zero PUBLIC ${DEPS})
# target_link_libraries(zebra_zero PUBLIC nmc)
find_package(fmt REQUIRED)
target_link_libraries(zebra_zero PRIVATE fmt::fmt)
target_link_libraries(zebra_zero PUBLIC rclcpp::rclcpp hardware_interface::hardware_interface controller_interface::controller_interface)

if(ZEBRA_ZERO_BUILD_REAL_HARDWARE)
  find_path(NMC_INCLUDE_DIR nmc/driver.h HINTS /home/bburns/src/nmc/include REQUIRED)
  find_library(NMC_LIBRARY newnmc HINTS /home/bburns/src/nmc/lib REQUIRED)
  include(cmake/NmcSerial.cmake)
  target_sources(zebra_zero PRIVATE src/real-hal.cpp)
  target_include_directories(zebra_zero PRIVATE "${NMC_INCLUDE_DIR}")
  target_link_libraries(zebra_zero PRIVATE "${NMC_LIBRARY}")
  zebra_zero_link_nmc_serial(zebra_zero "${NMC_LIBRARY}")
  target_compile_definitions(zebra_zero PRIVATE ZEBRA_ZERO_BUILD_REAL_HARDWARE)
endif()

find_package(rclcpp REQUIRED)
find_package(moveit_core REQUIRED)
find_package(Eigen3 REQUIRED)
add_library(zebra_zero_kinematics SHARED src/kinematics.cpp)
target_compile_features(zebra_zero_kinematics PRIVATE cxx_std_20)
target_link_libraries(zebra_zero_kinematics PRIVATE
  moveit_core::moveit_core pluginlib::pluginlib Eigen3::Eigen rclcpp::rclcpp)
pluginlib_export_plugin_description_file(moveit_core zebra_zero_kinematics.xml)
install(TARGETS zebra_zero_kinematics LIBRARY DESTINATION lib)

add_executable(zebra_zero_node
  src/zebra_zero_node.cpp)
target_link_libraries(zebra_zero_node PRIVATE rclcpp::rclcpp)

find_package(resource_retriever REQUIRED)
find_package(resource_retriever_service REQUIRED)
add_executable(robot_resource_server src/robot_resource_server.cpp)
target_compile_features(robot_resource_server PRIVATE cxx_std_17)
target_link_libraries(robot_resource_server PRIVATE
  rclcpp::rclcpp
  resource_retriever::resource_retriever
  resource_retriever_service::resource_retriever_service
)
#ament_target_dependencies(zebra_zero_node rclcpp)

# target_link_libraries(zebra_zero /home/bburns/src/libnmc/libnmc.a)

pluginlib_export_plugin_description_file(hardware_interface zebra_zero.xml)
pluginlib_export_plugin_description_file(controller_interface zebra_zero.xml)

install(TARGETS
  zebra_zero_node
  robot_resource_server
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
  find_package(srdfdom REQUIRED)
  find_package(urdf REQUIRED)
  find_program(XACRO_EXECUTABLE xacro REQUIRED)
  add_custom_command(
    OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/arm.urdf
    COMMAND ${XACRO_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/urdf/arm.urdf.xacro
      -o ${CMAKE_CURRENT_BINARY_DIR}/arm.urdf
    DEPENDS urdf/arm.urdf.xacro
    VERBATIM)
  ament_add_gtest(test_kinematics test/test_kinematics.cpp ${CMAKE_CURRENT_BINARY_DIR}/arm.urdf)
  target_compile_definitions(test_kinematics PRIVATE ARM_URDF="${CMAKE_CURRENT_BINARY_DIR}/arm.urdf")
  target_link_libraries(test_kinematics moveit_core::moveit_core pluginlib::pluginlib
    srdfdom::srdfdom urdf::urdf rclcpp::rclcpp)

  ament_add_gtest(test_hardware test/test_hardware.cpp)
  add_library(zebra_zero_test SHARED ${ZEBRA_ZERO_SOURCES})
  target_link_libraries(zebra_zero_test PRIVATE fmt::fmt)
  target_link_libraries(zebra_zero_test PUBLIC
    rclcpp::rclcpp
    hardware_interface::hardware_interface
    controller_interface::controller_interface
  )
  target_compile_definitions(zebra_zero_test PRIVATE ZEBRA_ZERO_SIMULATION_ONLY)
  target_compile_definitions(test_hardware PRIVATE ZEBRA_ZERO_SIMULATION_ONLY)
  target_link_libraries(test_hardware zebra_zero_test)

  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  # Avoid linting generated CMake files under the colcon install directory.
  find_package(ament_cmake_lint_cmake REQUIRED)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_lint_cmake)
  ament_lint_cmake(CMakeLists.txt cmake)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_targets(zebra_zero HAS_LIBRARY_TARGET)
ament_export_dependencies(${DEPS})
ament_package()
