cmake_minimum_required(VERSION 3.16)
project(modelidar LANGUAGES CXX)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# set the same behavior for windows as it is on linux
set(CMAKE_WINDOWS_EXPORT_ALL_SYMBOLS ON)

# find dependencies
set(THIS_PACKAGE_INCLUDE_DEPENDS
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

# Specify the required version of ros2_control
find_package(controller_manager 4.0.0)
# Handle the case where the required version is not found
if(NOT controller_manager_FOUND)
  message(FATAL_ERROR "ros2_control version 4.0.0 or higher is required. "
  "Are you using the correct branch of the ros2_control_demos repository?")
endif()

# find dependencies
find_package(backward_ros REQUIRED)
find_package(ament_cmake REQUIRED)
foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()
find_package(cxx-serial REQUIRED)

## COMPILE
add_library(
  modelidar
  SHARED
  hardware/modelidar_system.cpp
)

# PUBLIC: the public header modelidar_comms.hpp includes serial.h
target_link_libraries(modelidar PUBLIC cxx-serial)

target_compile_features(modelidar PUBLIC cxx_std_17)
target_include_directories(modelidar PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/hardware/include>
  $<INSTALL_INTERFACE:include/modelidar>
)
ament_target_dependencies(
  modelidar PUBLIC
  ${THIS_PACKAGE_INCLUDE_DEPENDS}
)

# /robot_pose from TF (launch/navigation.launch.py): ros2 run modelidar robot_pose_publisher
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
add_executable(robot_pose_publisher src/robot_pose_publisher.cpp)
target_compile_features(robot_pose_publisher PRIVATE cxx_std_17)
ament_target_dependencies(robot_pose_publisher rclcpp geometry_msgs tf2_ros)
install(TARGETS robot_pose_publisher DESTINATION lib/${PROJECT_NAME})

# Export hardware plugins
pluginlib_export_plugin_description_file(hardware_interface modelidar.xml)

# INSTALL
install(
  DIRECTORY hardware/include/
  DESTINATION include/modelidar
)
install(
  DIRECTORY launch urdf meshes worlds
  DESTINATION share/modelidar
)
install(
  DIRECTORY config udev
  DESTINATION share/modelidar
)
# Python nodes, installed without their .py extension. With colcon --symlink-install (the
# Docker image), a symlink to the source: install(PROGRAMS ... RENAME) would copy them, and a
# change would need a rebuild of the image instead of a restart of the container (the
# containers mount the source at the same path).
function(install_python_node source name)
  if(AMENT_CMAKE_SYMLINK_INSTALL)
    install(CODE "
      set(dir \"\$ENV{DESTDIR}\${CMAKE_INSTALL_PREFIX}/lib/${PROJECT_NAME}\")
      file(MAKE_DIRECTORY \"\${dir}\")
      file(CREATE_LINK \"${CMAKE_CURRENT_SOURCE_DIR}/${source}\" \"\${dir}/${name}\" SYMBOLIC)
    ")
  else()
    install(PROGRAMS ${source} DESTINATION lib/${PROJECT_NAME} RENAME ${name})
  endif()
endfunction()
# Fake robot motion for RViz (launch/demo_launch.py): ros2 run modelidar state_publisher
install_python_node(modelidar/mock_state_publisher.py state_publisher)
# Activates the board and the controllers once the board is there (launch/modelidar.launch.py)
install_python_node(modelidar/board_supervisor.py board_supervisor)
# Hard iron calibration of the magnetometer: ros2 run modelidar calibrate_magnetometer
install_python_node(modelidar/calibrate_magnetometer.py calibrate_magnetometer)
# Navigation (launch/navigation.launch.py): frontier exploration, waypoints for rosbridge
install_python_node(modelidar/explore.py explore)
install_python_node(modelidar/waypoint_bridge.py waypoint_bridge)
# /diagnostics and /robot_mode for status displays (launch/modelidar.launch.py)
install_python_node(modelidar/robot_status.py robot_status)
# Simulated lidar for tests on the PC (docs/developpement.md): ros2 run modelidar fake_lidar
install_python_node(modelidar/fake_lidar.py fake_lidar)


install(TARGETS modelidar
  EXPORT export_modelidar
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  # Serial protocol and wheel conversions, without hardware
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_modelidar_comms test/test_modelidar_comms.cpp)
  target_include_directories(test_modelidar_comms PRIVATE hardware/include)
  target_link_libraries(test_modelidar_comms cxx-serial)
  ament_target_dependencies(test_modelidar_comms hardware_interface)
endif()

## EXPORTS
ament_export_targets(export_modelidar HAS_LIBRARY_TARGET)
ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS} cxx-serial)
ament_package()