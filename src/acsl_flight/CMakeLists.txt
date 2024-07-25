cmake_minimum_required(VERSION 3.8)
project(acsl_flight)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(Boost 1.86 REQUIRED COMPONENTS log log_setup system filesystem thread)   # Most systems have 1.71.0. Change it to that if needed.

# include directories
include_directories(${Boost_INCLUDE_DIRS}
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/utils/json/include/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/utils/eigen/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/flight_main/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/flight_bridge/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/read_pix/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/vehicle_class/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/control/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/mocap/io_context/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/mocap/udp_driver/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/mocap/udp_socket/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/mocap/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/utils/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/utils/flight_log/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/utils/lyapunov_solver/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/utils/control_algorithm_base/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/flight_params/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/utils/user_defined_trajectory_base/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/piecewise_polynomial_trajectory/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/control/platforms/qrbp/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/control/platforms/qrbp/control_algorithms/PID/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/control/platforms/qrbp/control_algorithms/MRAC_PID/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/control/platforms/qrbp/control_algorithms/PID_OMEGA/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/control/platforms/rostestdrone/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/control/platforms/rostestdrone/control_algorithms/PID/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/control/platforms/rostestdrone/control_algorithms/MRAC_PID/)

# add source files
set(SOURCES
  src/flight_main/flight_main.cpp
  src/flight_bridge/flight_bridge.cpp
  src/read_pix/read_pix.cpp
  src/control/control.cpp
  src/vehicle_class/vehicle_class.cpp
  src/mocap/io_context/io_context.cpp
  src/mocap/udp_driver/udp_driver.cpp
  src/mocap/udp_socket/udp_socket.cpp
  src/mocap/mocap.cpp
  src/flight_params/flight_params.cpp
  src/piecewise_polynomial_trajectory/piecewise_polynomial_trajectory.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/include/utils/lyapunov_solver/continuous_lyapunov_equation.cpp
  src/control/platforms/qrbp/control_algorithms/PID/PID.cpp
  src/control/platforms/qrbp/control_algorithms/PID/PID_logger.cpp
  src/control/platforms/qrbp/control_algorithms/PID_OMEGA/PID_OMEGA.cpp
  src/control/platforms/qrbp/control_algorithms/PID_OMEGA/PID_OMEGA_logger.cpp
  src/control/platforms/qrbp/control_algorithms/MRAC_PID/MRAC_PID.cpp
  src/control/platforms/qrbp/control_algorithms/MRAC_PID/MRAC_PID_logger.cpp
  src/control/platforms/rostestdrone/control_algorithms/PID/PID_TD.cpp
  src/control/platforms/rostestdrone/control_algorithms/PID/PID_TD_logger.cpp
  src/control/platforms/rostestdrone/control_algorithms/MRAC_PID/MRAC_PID_TD.cpp
  src/control/platforms/rostestdrone/control_algorithms/MRAC_PID/MRAC_PID_TD_logger.cpp
  )

# add executable
add_executable(start ${SOURCES})

# Link against Boost libraries
target_link_libraries(start ${Boost_LIBRARIES})

# ament dependencies
ament_target_dependencies(start rclcpp px4_msgs std_msgs lifecycle_msgs rclcpp_lifecycle)

# install targets
install(TARGETS
  start
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # uncomment the line when a copyright and license is not present in all source files
  #set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # uncomment the line when this package is not in a git repo
  #set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

# export ament dependencies
ament_export_dependencies(rclcpp px4_msgs std_msgs lifecycle_msgs)

ament_package()
