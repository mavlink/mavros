cmake_minimum_required(VERSION 3.10)
project(test_mavros)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  ${PROJECT_NAME}/apm_sitl.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME apm_sitl
)

if(BUILD_TESTING)
  # NOTE(vooon): Does not support our custom triple-license, tiered to make it to work.
  list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_copyright)

  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  # Flies a simulated ArduCopter. Skipped unless MAVROS_TEST_SITL=1: it downloads
  # the pinned autopilot binary.
  ament_add_pytest_test(apm_copter test/test_apm_copter.py
    TIMEOUT 600
  )
endif()

ament_package()
