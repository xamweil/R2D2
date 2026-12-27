cmake_minimum_required(VERSION 3.8)
project(motor_control
  VERSION 0.1
  LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(serial_msg REQUIRED)
find_package(tcp_msg REQUIRED)
find_package(leg_msg REQUIRED)

# include(FetchContent)
# FetchContent_Declare(
#   serial
#   GIT_REPOSITORY https://github.com/RoverRobotics-forks/serial-ros2.git
#   GIT_TAG        ae46504ae7d4a199ea9bba0e73a6f083bf172f80
# )
# FetchContent_MakeAvailable(serial)

add_executable(${PROJECT_NAME}
  src/main.cpp
  src/MotorControl.cpp
  src/SerialPort.cpp
)

ament_target_dependencies(${PROJECT_NAME} rclcpp serial_msg tcp_msg leg_msg)
# target_link_libraries(${PROJECT_NAME} serial)
#
# target_include_directories(${PROJECT_NAME} PRIVATE
#   $<BUILD_INTERFACE:${serial_SOURCE_DIR}/include>
# )

install(TARGETS
  ${PROJECT_NAME} 
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}/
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
endif()

ament_package()
