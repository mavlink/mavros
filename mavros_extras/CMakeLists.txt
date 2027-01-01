cmake_minimum_required(VERSION 3.10)
project(mavros_extras)

# Default to C++20
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
  #set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++2a")
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  # we dont use add_compile_options with pedantic in message packages
  # because the Python C extensions dont comply with it
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -Wextra -Wpedantic")
endif()
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wcomment")

# Allow GNU extensions (-std=gnu++20)
set(CMAKE_C_EXTENSIONS ON)
set(CMAKE_CXX_EXTENSIONS ON)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# find mavros dependencies
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rcpputils REQUIRED)
find_package(message_filters REQUIRED)

find_package(mavlink REQUIRED)
find_package(mavros REQUIRED)
find_package(libmavconn REQUIRED)

find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)

## Find GeographicLib
# Append to CMAKE_MODULE_PATH since debian/ubuntu installs
# FindGeographicLib.cmake in a nonstand location
set(CMAKE_MODULE_PATH "${CMAKE_MODULE_PATH};/usr/share/cmake/geographiclib")
find_package(GeographicLib REQUIRED)

find_package(angles REQUIRED)
find_package(eigen_stl_containers REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(urdf REQUIRED)

find_package(diagnostic_msgs REQUIRED)
find_package(diagnostic_updater REQUIRED)

find_package(geographic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

include_directories(
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

include_directories(
  ${mavlink_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  ${GeographicLib_INCLUDE_DIRS}
  ${libmavconn_INCLUDE_DIRS}
  ${mavros_INCLUDE_DIRS}
)

if(rclcpp_VERSION VERSION_LESS 9.0.0)
  add_definitions(
    -DUSE_OLD_DECLARE_PARAMETER
  )
endif()

if(rclcpp_VERSION VERSION_LESS 17.0.0)
  # Humble and older
  add_definitions(
    -DUSE_OLD_RMW_QOS
    -DUSE_OLD_TF2_ROS
  )
endif()

if(message_filters_VERSION VERSION_LESS 5.0.0)
  # Jazzy and older
  add_definitions(
    -DUSE_OLD_RMW_QOS_MESSAGE_FILTERS
  )
endif()

# [[[cog:
# import mavros_cog
# ]]]
# [[[end]]] (sum: 1B2M2Y8Asg)

add_library(mavros_extras_plugins SHARED
  # [[[cog:
  # mavros_cog.outl_glob_files('src/plugins')
  # ]]]
  src/plugins/3dr_radio.cpp
  src/plugins/adsb.cpp
  src/plugins/cam_imu_sync.cpp
  src/plugins/camera.cpp
  src/plugins/cellular_status.cpp
  src/plugins/companion_process_status.cpp
  src/plugins/debug_value.cpp
  src/plugins/distance_sensor.cpp
  src/plugins/esc_status.cpp
  src/plugins/esc_telemetry.cpp
  src/plugins/fake_gps.cpp
  src/plugins/gimbal_control.cpp
  src/plugins/gps_input.cpp
  src/plugins/gps_rtk.cpp
  src/plugins/gps_status.cpp
  src/plugins/guided_target.cpp
  src/plugins/hil.cpp
  src/plugins/landing_target.cpp
  src/plugins/log_transfer.cpp
  src/plugins/mag_calibration_status.cpp
  src/plugins/mocap_pose_estimate.cpp
  src/plugins/mount_control.cpp
  src/plugins/obstacle_distance.cpp
  src/plugins/obstacle_distance_3d.cpp
  src/plugins/odom.cpp
  src/plugins/onboard_computer_status.cpp
  src/plugins/open_drone_id.cpp
  src/plugins/optical_flow.cpp
  src/plugins/play_tune.cpp
  src/plugins/px4flow.cpp
  src/plugins/rangefinder.cpp
  src/plugins/sim_state.cpp
  src/plugins/terrain.cpp
  src/plugins/trajectory.cpp
  src/plugins/tunnel.cpp
  src/plugins/vfr_hud.cpp
  src/plugins/vibration.cpp
  src/plugins/vision_pose_estimate.cpp
  src/plugins/vision_speed_estimate.cpp
  src/plugins/wheel_odometry.cpp
  # [[[end]]] (sum: E3zv4+Yl1z)
)
target_link_libraries(mavros_extras_plugins PUBLIC
  ${geographic_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${mavros_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${std_srvs_TARGETS}
  ${trajectory_msgs_TARGETS}
  ${diagnostic_msgs_TARGETS}
  angles::angles
  diagnostic_updater::diagnostic_updater
  geographic_msgs::validation
  message_filters::message_filters
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_components::component
  rclcpp_components::component_manager
  rcpputils::rcpputils
  sensor_msgs::sensor_msgs_library
  tf2_eigen::tf2_eigen
  tf2_ros::static_transform_broadcaster_node
  tf2_ros::tf2_ros
  ${mavros_LIBRARIES}
)
pluginlib_export_plugin_description_file(mavros mavros_plugins.xml)

add_library(mavros_extras SHARED
  # [[[cog:
  # mavros_cog.outl_glob_files('src/lib')
  # ]]]
  src/lib/servo_state_publisher.cpp
  # [[[end]]] (sum: o85DxxxWf2)
)
target_link_libraries(mavros_extras PUBLIC
  ${mavros_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  rclcpp::rclcpp
  rclcpp_components::component
  rclcpp_components::component_manager
  sensor_msgs::sensor_msgs_library
  urdf::urdf
  ${mavros_LIBRARIES}
)
rclcpp_components_register_node(mavros_extras PLUGIN "mavros::extras::ServoStatePublisher" EXECUTABLE servo_state_publisher)

# yaml-cpp is required for Jazzy and newer
if(rclcpp_VERSION VERSION_GREATER_EQUAL 22.0.0)
  find_package(yaml-cpp REQUIRED)
  target_link_libraries(mavros_extras_plugins PUBLIC yaml-cpp::yaml-cpp)
  target_link_libraries(mavros_extras PUBLIC yaml-cpp::yaml-cpp)
else()
  find_package(yaml_cpp_vendor REQUIRED)
  target_link_libraries(mavros_extras_plugins PUBLIC yaml-cpp)
  target_link_libraries(mavros_extras PUBLIC yaml-cpp)
endif()

install(TARGETS mavros_extras mavros_extras_plugins
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

# Python terrain server library + entry-point
ament_python_install_package(${PROJECT_NAME}
  SETUP_CFG setup.cfg
)
install(PROGRAMS
  scripts/terrain_server
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_gmock REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  find_package(ament_lint_auto REQUIRED)

  # NOTE(vooon): Does not support our custom triple-license, tiered to make it to work.
  list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_copyright)

  # Old releases has different uncrustify config, disable for < Jazzy
  if(rclcpp_VERSION VERSION_LESS 22.0.0)
    list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_uncrustify)
  endif()

  ament_lint_auto_find_test_dependencies()

  ament_add_pytest_test(test_srtm test/test_srtm.py)

  # Plugin tests reuse the TestUAS fixture from mavros/test, so they need the
  # mavros source tree next to this package (as in this repository).
  set(MAVROS_TEST_HELPERS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../mavros/test")
  if(EXISTS "${MAVROS_TEST_HELPERS_DIR}/test_plugin_helpers.hpp")
    function(mavros_extras_add_plugin_test name source)
      ament_add_gtest(${name} ${source})
      target_include_directories(${name} PRIVATE ${MAVROS_TEST_HELPERS_DIR})
      target_link_libraries(${name}
        ${geometry_msgs_TARGETS}
        ${mavros_msgs_TARGETS}
        ${nav_msgs_TARGETS}
        ${sensor_msgs_TARGETS}
        ${std_msgs_TARGETS}
        diagnostic_updater::diagnostic_updater
        message_filters::message_filters
        pluginlib::pluginlib
        rclcpp::rclcpp
        rcpputils::rcpputils
        tf2_eigen::tf2_eigen
        tf2_ros::tf2_ros
        ${mavros_LIBRARIES}
        ${libmavconn_LIBRARIES}
        ${GeographicLib_LIBRARIES}
      )
    endfunction()

    mavros_extras_add_plugin_test(mavros-extras-plugin-wheel-odometry
      test/test_wheel_odometry.cpp)
    mavros_extras_add_plugin_test(mavros-extras-plugin-wheel-odometry-twist
      test/test_wheel_odometry_twist.cpp)
    mavros_extras_add_plugin_test(mavros-extras-plugin-rangefinder-frame
      test/test_rangefinder_frame.cpp)
    mavros_extras_add_plugin_test(mavros-extras-plugin-optical-flow test/test_optical_flow.cpp)
    mavros_extras_add_plugin_test(mavros-extras-plugin-vision-pose
      test/test_vision_pose_estimate.cpp)
    mavros_extras_add_plugin_test(mavros-extras-plugin-vision-speed
      test/test_vision_speed_estimate.cpp)
    mavros_extras_add_plugin_test(mavros-extras-plugin-landing-target
      test/test_landing_target.cpp)
    mavros_extras_add_plugin_test(mavros-extras-plugin-gps-rtk-timestamp
      test/test_gps_rtk_timestamp.cpp)
    mavros_extras_add_plugin_test(mavros-extras-plugin-sim-state-frames
      test/test_sim_state_frames.cpp)
    mavros_extras_add_plugin_test(mavros-extras-plugin-guided-target
      test/test_guided_target.cpp)
    mavros_extras_add_plugin_test(mavros-extras-plugin-esc-status test/test_esc_status.cpp)
    mavros_extras_add_plugin_test(mavros-extras-plugin-mount-control
      test/test_mount_control.cpp)
    mavros_extras_add_plugin_test(mavros-extras-plugin-debug-value
      test/test_debug_value.cpp)
    mavros_extras_add_plugin_test(mavros-extras-plugin-gimbal-control
      test/test_gimbal_control.cpp)
    mavros_extras_add_plugin_test(mavros-extras-plugin-distance-sensor
      test/test_distance_sensor.cpp)
    if(rclcpp_VERSION VERSION_GREATER_EQUAL 22.0.0)
      target_link_libraries(mavros-extras-plugin-distance-sensor yaml-cpp::yaml-cpp)
    else()
      target_link_libraries(mavros-extras-plugin-distance-sensor yaml-cpp)
    endif()
  else()
    message(STATUS "mavros test helpers not found, skipping mavros_extras plugin tests")
  endif()
endif()

#ament_export_dependencies(console_bridge)
ament_export_include_directories(include)
ament_export_libraries(mavros_extras)
ament_export_dependencies(eigen3_cmake_module)
ament_export_dependencies(Eigen3)
#ament_export_targets(mavros_node)
ament_package()

# vim: ts=2 sw=2 et:
