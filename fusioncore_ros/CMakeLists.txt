cmake_minimum_required(VERSION 3.16)
project(fusioncore_ros VERSION 0.5.1)

# Default to Release when the caller has not chosen. A plain "colcon build" sets
# no build type, which means no optimisation flags at all, and Eigen without
# inlining is drastically slower: the consistency suite took 298 s that way and
# 4.3 s at -O3, a factor of 69. That is the difference between a 23-state UKF
# holding 100 Hz on a Raspberry Pi and starving. An explicit -DCMAKE_BUILD_TYPE
# still wins, so debug builds are unaffected.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

# Non-ROS deps not picked up by ament_auto_find_build_dependencies()
find_package(Eigen3 REQUIRED)
find_package(PROJ QUIET)
if(NOT PROJ_FOUND)
  # PROJ 8 (Ubuntu 22.04 / Humble) ships no CMake config; fall back to pkg-config
  find_package(PkgConfig REQUIRED)
  pkg_check_modules(PROJ REQUIRED proj)
  if(NOT TARGET PROJ::proj)
    add_library(PROJ::proj INTERFACE IMPORTED)
    target_include_directories(PROJ::proj INTERFACE ${PROJ_INCLUDE_DIRS})
    target_link_libraries(PROJ::proj INTERFACE ${PROJ_LINK_LIBRARIES})
  endif()
endif()

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/FromLL.srv"
  "msg/GnssStatus.msg"
  "msg/FilterHealth.msg"
  DEPENDENCIES geographic_msgs geometry_msgs std_msgs
)

ament_auto_add_executable(fusioncore_node
  src/fusion_node.cpp
)

rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(fusioncore_node
  ${cpp_typesupport_target}
  Eigen3::Eigen
  PROJ::proj
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_proj_axis_order tests/test_proj_axis_order.cpp)
  target_link_libraries(test_proj_axis_order PROJ::proj)

  ament_add_gtest(test_imu_orientation_validity tests/test_imu_orientation_validity.cpp)

  ament_add_gtest(test_stale_rate tests/test_stale_rate.cpp)
  target_include_directories(test_stale_rate PRIVATE include)

  ament_add_gtest(test_gnss_dop_gate_warning tests/test_gnss_dop_gate_warning.cpp)
  target_include_directories(test_gnss_dop_gate_warning PRIVATE include)

  ament_add_gtest(test_min_satellites_gate tests/test_min_satellites_gate.cpp)
  target_include_directories(test_min_satellites_gate PRIVATE include)

  ament_add_gtest(test_gnss_frame tests/test_gnss_frame.cpp)
  ament_add_gtest(test_lever_arm_config tests/test_lever_arm_config.cpp)
  target_include_directories(test_lever_arm_config PRIVATE include)
  target_include_directories(test_gnss_frame PRIVATE include)

  # Launches the real node and asserts /fromLL is advertised with the type
  # nav2_waypoint_follower binds. A different-but-identical type is invisible to
  # Nav2 and only a real typed client catches it, which is how issue #73 shipped
  # from v0.2.1 through 0.3.4 with nothing complaining.
  find_package(launch_testing_ament_cmake QUIET)
  if(launch_testing_ament_cmake_FOUND)
    add_launch_test(tests/test_from_ll_service.py TIMEOUT 180)
    add_launch_test(tests/test_rl_interface_conformance.py TIMEOUT 180)
    add_launch_test(tests/test_gnss_lever_arm_tf.py TIMEOUT 180)
    add_launch_test(tests/test_sensor_wait_order.py TIMEOUT 180)
  else()
    message(WARNING "launch_testing_ament_cmake not found: skipping the /fromLL service type test")
  endif()

  # Starts the real node and reads back resolved parameters, because a profile that
  # only looks right in the source is the PR #129 failure mode: the layering has to
  # be checked against what rcl actually resolved, not against what the code intends.
  find_package(ament_cmake_pytest QUIET)
  if(ament_cmake_pytest_FOUND)
    ament_add_pytest_test(test_platform_profile tests/test_platform_profile.py TIMEOUT 600)
  else()
    message(WARNING "ament_cmake_pytest not found: skipping the platform profile test")
  endif()
endif()

ament_auto_package()
