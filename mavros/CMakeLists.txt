cmake_minimum_required(VERSION 3.10)
project(mavros)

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
find_package(rcl REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rcpputils REQUIRED)
find_package(message_filters REQUIRED)

find_package(mavlink REQUIRED)
find_package(libmavconn REQUIRED)
find_package(console_bridge REQUIRED)
#find_package(rosconsole_bridge REQUIRED)  # XXX TODO: connect libmavconn loggers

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

find_package(diagnostic_msgs REQUIRED)
find_package(diagnostic_updater REQUIRED)

find_package(geographic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)

include_directories(
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

include_directories(
  ${mavlink_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  ${GeographicLib_INCLUDE_DIRS}
  ${libmavconn_INCLUDE_DIRS}
)

## Check if the datasets are installed
include(CheckGeographicLibDatasets)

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

add_library(mavros SHARED
  # [[[cog:
  # mavros_cog.outl_glob_files('src/lib')
  # ]]]
  src/lib/enum_sensor_orientation.cpp
  src/lib/enum_to_string.cpp
  src/lib/ftf_frame_conversions.cpp
  src/lib/ftf_quaternion_utils.cpp
  src/lib/mavros_router.cpp
  src/lib/mavros_uas.cpp
  src/lib/plugin.cpp
  src/lib/uas_ap.cpp
  src/lib/uas_data.cpp
  src/lib/uas_executor.cpp
  src/lib/uas_stringify.cpp
  src/lib/uas_tf.cpp
  src/lib/uas_timesync.cpp
  # [[[end]]] (sum: MjnRb8h5gp)
)
target_link_libraries(mavros PUBLIC
  ${mavros_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${diagnostic_msgs_TARGETS}
  ${tf2_msgs_TARGETS}
  diagnostic_updater::diagnostic_updater
  pluginlib::pluginlib
  rcl::rcl
  rclcpp::rclcpp
  rclcpp_components::component
  rclcpp_components::component_manager
  rcpputils::rcpputils
  sensor_msgs::sensor_msgs_library
  tf2_eigen::tf2_eigen
  tf2_ros::static_transform_broadcaster_node
  tf2_ros::tf2_ros
  ${libmavconn_LIBRARIES}
  ${GeographicLib_LIBRARIES}
)
rclcpp_components_register_nodes(mavros "mavros::router::Router" "mavros::uas::UAS")

add_library(mavros_plugins SHARED
  # [[[cog:
  # mavros_cog.outl_glob_files('src/plugins')
  # ]]]
  src/plugins/actuator_control.cpp
  src/plugins/altitude.cpp
  src/plugins/command.cpp
  src/plugins/dummy.cpp
  src/plugins/ftp.cpp
  src/plugins/geofence.cpp
  src/plugins/global_position.cpp
  src/plugins/home_position.cpp
  src/plugins/imu.cpp
  src/plugins/local_position.cpp
  src/plugins/manual_control.cpp
  src/plugins/mission_protocol_base.cpp
  src/plugins/nav_controller_output.cpp
  src/plugins/param.cpp
  src/plugins/rallypoint.cpp
  src/plugins/rc_io.cpp
  src/plugins/setpoint_accel.cpp
  src/plugins/setpoint_attitude.cpp
  src/plugins/setpoint_position.cpp
  src/plugins/setpoint_raw.cpp
  src/plugins/setpoint_trajectory.cpp
  src/plugins/setpoint_velocity.cpp
  src/plugins/sys_status.cpp
  src/plugins/sys_time.cpp
  src/plugins/waypoint.cpp
  src/plugins/wind_estimation.cpp
  # [[[end]]] (sum: zPVsGlbp3M)
)
add_dependencies(mavros_plugins
  mavros
)
target_link_libraries(mavros_plugins PUBLIC
  mavros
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
)
pluginlib_export_plugin_description_file(mavros mavros_plugins.xml)

add_executable(mavros_node src/mavros_node.cpp)
target_link_libraries(mavros_node mavros)

ament_python_install_package(${PROJECT_NAME})

# NOTE(vooon): for some reason console_scripts do not work with ament_python!
install(PROGRAMS scripts/mav
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS mavros mavros_node mavros_plugins
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS scripts/install_geographiclib_datasets.sh
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_gmock REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  # NOTE(vooon): explicit call to find dependencies for ament_lint
  # ament_find_gtest()
  # ament_find_gmock()

  # NOTE(vooon): without that cppcheck fails on tests cpp files
  # list(APPEND ament_cmake_cppcheck_ADDITIONAL_INCLUDE_DIRS "${GMOCK_INCLUDE_DIRS}")
  # list(APPEND ament_cmake_cppcheck_ADDITIONAL_INCLUDE_DIRS "${GTEST_INCLUDE_DIRS}")
  # list(APPEND ament_cmake_cppcheck_ADDITIONAL_INCLUDE_DIRS "${EIGEN3_INCLUDE_DIRS}")
  # set(ament_cmake_cppcheck_LANGUAGE "c++")

  # NOTE(vooon): i prefer black style, which uses double quotes
  set(ament_cmake_flake8_CONFIG_FILE "./setup.cfg")

  # NOTE(vooon): tired to provide more and more macro
  list(APPEND ament_cmake_cppcheck_ADDITIONAL_EXCLUDE "./test/*.cpp")

  # NOTE(vooon): cpplint complains about generated lines too long. Nothing more.
  # XXX(vooon): don't work for Foxy!
  # list(APPEND ament_cmake_cpplint_ADDITIONAL_EXCLUDE "./src/lib/enum_to_string.cpp")

  find_package(ament_lint_auto REQUIRED)

  # NOTE(vooon): Does not support our custom triple-license, tiered to make it to work.
  list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_copyright)

  # Old releases has different uncrustify config, disable for < Jazzy
  if(rclcpp_VERSION VERSION_LESS 22.0.0)
    list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_uncrustify)
  endif()

  ament_lint_auto_find_test_dependencies()

  ament_add_gtest(libmavros-frame-conversions-test test/test_frame_conversions.cpp)
  target_link_libraries(libmavros-frame-conversions-test mavros)

  ament_add_gtest(libmavros-sensor-orientation-test test/test_sensor_orientation.cpp)
  target_link_libraries(libmavros-sensor-orientation-test mavros)

  ament_add_gtest(libmavros-quaternion-utils-test test/test_quaternion_utils.cpp)
  target_link_libraries(libmavros-quaternion-utils-test mavros)

  ament_add_gmock(mavros-router-test test/test_router.cpp)
  target_link_libraries(mavros-router-test
    mavros
    ${mavros_msgs_TARGETS}
  )

  find_package(ament_cmake_google_benchmark REQUIRED)
  ament_add_gtest(mavros-router-e2e test/test_router_e2e.cpp)
  target_link_libraries(mavros-router-e2e
    mavros
    ${mavros_msgs_TARGETS}
  )

  ament_add_google_benchmark_executable(mavros-router-benchmark test/test_router_benchmark.cpp)
  target_link_libraries(mavros-router-benchmark
    mavros
    ${mavros_msgs_TARGETS}
  )
  ament_add_google_benchmark_test(mavros-router-benchmark
    TIMEOUT 120
  )

  ament_add_google_benchmark_executable(mavros-router-select-benchmark test/test_router_select_benchmark.cpp)
  target_link_libraries(mavros-router-select-benchmark
    mavros
    ${mavros_msgs_TARGETS}
  )
  ament_add_google_benchmark_test(mavros-router-select-benchmark
    TIMEOUT 120
  )

  # Link-to-link forwarding (UDP in, route, UDP out). Not registered as a
  # test: run it manually to compare builds.
  ament_add_google_benchmark_executable(mavros-router-forward-benchmark test/test_router_forward_benchmark.cpp)
  target_link_libraries(mavros-router-forward-benchmark
    mavros
    ${mavros_msgs_TARGETS}
  )

  ament_add_gmock(mavros-uas-test test/test_uas.cpp)
  target_link_libraries(mavros-uas-test
    mavros
    ${mavros_msgs_TARGETS}
  )

  ament_add_gtest(mavros-plugin-mission test/test_mission_flow.cpp)
  target_link_libraries(mavros-plugin-mission
    mavros
    ${mavros_msgs_TARGETS}
  )

  ament_add_gtest(mavros-plugin-param test/test_param.cpp)
  target_link_libraries(mavros-plugin-param
    mavros
    ${mavros_msgs_TARGETS}
  )

  ament_add_gtest(mavros-plugin-setpoint-trajectory test/test_setpoint_trajectory.cpp)
  target_link_libraries(mavros-plugin-setpoint-trajectory
    mavros ${nav_msgs_TARGETS} ${std_srvs_TARGETS} ${trajectory_msgs_TARGETS}
  )

  ament_add_gtest(mavros-plugin-setpoint-attitude-body-rate
    test/test_setpoint_attitude_body_rate.cpp)
  target_link_libraries(mavros-plugin-setpoint-attitude-body-rate
    mavros
    ${geometry_msgs_TARGETS}
    ${mavros_msgs_TARGETS}
  )

  ament_add_gtest(mavros-plugin-command test/test_command.cpp)
  target_link_libraries(mavros-plugin-command
    mavros
    ${mavros_msgs_TARGETS}
  )

  ament_add_gtest(mavros-plugin-sys-status test/test_sys_status.cpp)
  target_link_libraries(mavros-plugin-sys-status
    mavros
    ${mavros_msgs_TARGETS}
  )

  ament_add_gtest(mavros-plugin-battery-unknown test/test_battery_unknown.cpp)
  target_link_libraries(mavros-plugin-battery-unknown
    mavros
    ${mavros_msgs_TARGETS}
    ${sensor_msgs_TARGETS}
  )

  ament_add_gtest(mavros-plugin-attitude-covariance test/test_attitude_covariance.cpp)
  target_link_libraries(mavros-plugin-attitude-covariance
    mavros
    ${geometry_msgs_TARGETS}
    ${mavros_msgs_TARGETS}
    ${nav_msgs_TARGETS}
    ${sensor_msgs_TARGETS}
  )

  ament_add_gtest(mavros-plugin-source-selection test/test_source_selection.cpp)
  target_link_libraries(mavros-plugin-source-selection
    mavros
    ${geometry_msgs_TARGETS}
    ${mavros_msgs_TARGETS}
    ${sensor_msgs_TARGETS}
  )

  ament_add_gtest(mavros-plugin-imu-mag test/test_imu_mag.cpp)
  target_link_libraries(mavros-plugin-imu-mag
    mavros
    ${mavros_msgs_TARGETS}
    ${sensor_msgs_TARGETS}
  )

  ament_add_gtest(mavros-plugin-local-position-cov test/test_local_position_covariance.cpp)
  target_link_libraries(mavros-plugin-local-position-cov
    mavros
    ${geometry_msgs_TARGETS}
    ${mavros_msgs_TARGETS}
    ${nav_msgs_TARGETS}
    ${sensor_msgs_TARGETS}
  )

  ament_add_gtest(mavros-plugin-global-position-cov test/test_global_position_covariance.cpp)
  target_link_libraries(mavros-plugin-global-position-cov
    mavros angles::angles
    ${geometry_msgs_TARGETS}
    ${nav_msgs_TARGETS}
    ${sensor_msgs_TARGETS}
  )

  ament_add_gtest(mavros-plugin-wind-estimation-cov test/test_wind_estimation_covariance.cpp)
  target_link_libraries(mavros-plugin-wind-estimation-cov
    mavros angles::angles
    ${geometry_msgs_TARGETS}
    ${sensor_msgs_TARGETS}
  )

  ament_add_gtest(mavros-plugin-home-position-frame test/test_home_position_frame.cpp)
  target_link_libraries(mavros-plugin-home-position-frame
    mavros
    ${geographic_msgs_TARGETS}
    ${geometry_msgs_TARGETS}
    ${mavros_msgs_TARGETS}
    ${std_srvs_TARGETS}
  )

  ament_add_gtest(mavros-plugin-setpoint-global-altitude test/test_setpoint_global_altitude.cpp)
  target_link_libraries(mavros-plugin-setpoint-global-altitude
    mavros
    ${geographic_msgs_TARGETS}
    ${geometry_msgs_TARGETS}
    ${mavros_msgs_TARGETS}
  )

  ament_add_gtest(mavros-plugin-sys-time test/test_sys_time.cpp)
  target_link_libraries(mavros-plugin-sys-time
    mavros
    ${mavros_msgs_TARGETS}
  )

  # Regression test for #2294: plugin sub-nodes must apply process params files.
  ament_add_gtest(mavros-plugin-params-test test/test_plugin_params.cpp)
  target_link_libraries(mavros-plugin-params-test
    mavros
    ${mavros_msgs_TARGETS}
  )
  target_compile_definitions(mavros-plugin-params-test PRIVATE
    TEST_PLUGIN_PARAMS_YAML="${CMAKE_CURRENT_SOURCE_DIR}/test/test_plugin_params.yaml"
  )

  # Regression test for #2323: FTP plugin alignment-safe header and data accessors.
  ament_add_gtest(mavros-ftp-test test/test_ftp.cpp)
  target_link_libraries(mavros-ftp-test
    mavros
    ${mavros_msgs_TARGETS}
    ${std_srvs_TARGETS}
  )

  ament_add_pytest_test(mavros_py_test test/mavros_py
    PYTHON_EXECUTABLE "${PYTHON_EXECUTABLE}"
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_BINARY_DIR}
  )
endif()

#ament_export_dependencies(console_bridge)
ament_export_include_directories(include)
ament_export_libraries(mavros)
ament_export_dependencies(eigen3_cmake_module)
ament_export_dependencies(Eigen3)
#ament_export_targets(mavros_node)
ament_package()

# vim: ts=2 sw=2 et:
