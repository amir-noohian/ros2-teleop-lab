cmake_minimum_required(VERSION 3.5)
project(teleop_nodes)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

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

add_executable(architecture_check src/architecture_check.cpp)

install(TARGETS architecture_check
  DESTINATION lib/${PROJECT_NAME}
)

find_package(rclcpp REQUIRED)

find_package(teleop_interfaces REQUIRED)

find_package(std_srvs REQUIRED)

find_package(rclcpp_action REQUIRED)

find_package(realtime_tools REQUIRED)

find_package(rcl_interfaces REQUIRED)

find_package(rclcpp_lifecycle REQUIRED)

add_executable(lifecycle_demo src/lifecycle_demo.cpp)
ament_target_dependencies(lifecycle_demo rclcpp rclcpp_lifecycle std_msgs)
install(TARGETS lifecycle_demo DESTINATION lib/${PROJECT_NAME})

add_executable(leader src/leader.cpp)
ament_target_dependencies(leader rclcpp std_msgs teleop_interfaces std_srvs)
install(TARGETS leader
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(follower src/follower.cpp)
ament_target_dependencies(follower
  rclcpp rclcpp_action std_msgs teleop_interfaces realtime_tools rcl_interfaces rclcpp_lifecycle)
install(TARGETS follower DESTINATION lib/${PROJECT_NAME})

add_executable(reset_leader src/reset_leader.cpp)
ament_target_dependencies(reset_leader rclcpp std_srvs)
install(TARGETS reset_leader DESTINATION lib/${PROJECT_NAME})

add_executable(collect_samples_client src/collect_samples_client.cpp)
ament_target_dependencies(collect_samples_client rclcpp rclcpp_action teleop_interfaces)
install(TARGETS collect_samples_client DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

add_executable(teleop_pair src/teleop_pair.cpp)
ament_target_dependencies(teleop_pair rclcpp teleop_interfaces)
install(TARGETS teleop_pair DESTINATION lib/${PROJECT_NAME})

add_executable(ros_rtt src/ros_rtt.cpp)
ament_target_dependencies(ros_rtt rclcpp teleop_interfaces)
install(TARGETS ros_rtt DESTINATION lib/${PROJECT_NAME})

add_executable(udp_echo src/udp_echo.cpp)
install(TARGETS udp_echo DESTINATION lib/${PROJECT_NAME})

find_package(Threads REQUIRED)
add_executable(udp_probe src/udp_probe.cpp)
target_link_libraries(udp_probe Threads::Threads)
install(TARGETS udp_probe DESTINATION lib/${PROJECT_NAME})


ament_package()
