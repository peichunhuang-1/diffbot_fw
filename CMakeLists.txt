cmake_minimum_required(VERSION 3.16)
project(diffbot_fw LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(fw REQUIRED)
find_package(sensor_msgs REQUIRED)    # the wheels' JointState (types/wheels_ros.hpp)
find_package(geometry_msgs REQUIRED)  # Twist, PoseStamped, TransformStamped
find_package(nav_msgs REQUIRED)       # Odometry
find_package(std_msgs REQUIRED)       # Bool (/estop)
find_package(std_srvs REQUIRED)       # Trigger (/reset_odom)

# Builds every block under algorithms/, devices/, types/ and params/ and writes the package's manifest
fw_add_blocks(LIBRARIES fw::ros fw::image ${sensor_msgs_TARGETS} ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS}
              ${std_msgs_TARGETS} ${std_srvs_TARGETS})

# The robot's description, so that an installed diffbot_fw also gives it (share/diffbot_fw/robots/diffbot)
install(DIRECTORY robots DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  # The wheel loop on the test world: step response, estop, go-to-goal (tests/check_wheel_loop.py)
  add_test(NAME wheel_loop COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/tests/check_wheel_loop.py
           --project ${CMAKE_CURRENT_SOURCE_DIR})
  set_tests_properties(wheel_loop PROPERTIES TIMEOUT 300)
endif()

ament_package()
