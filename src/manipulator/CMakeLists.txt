cmake_minimum_required(VERSION 3.8)
project(manipulator)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(control_msgs REQUIRED)

add_executable(controller src/manipulator_terminal.cpp)
ament_target_dependencies(controller
  rclcpp
  rclcpp_action
  trajectory_msgs
  control_msgs
)
add_executable(terminal src/terminal_reader.cpp)
ament_target_dependencies(terminal
  rclcpp
  rclcpp_action
  trajectory_msgs
  control_msgs
)
add_executable(commander src/manipulator_commander.cpp)
ament_target_dependencies(commander
  rclcpp
  rclcpp_action
  trajectory_msgs
  control_msgs
)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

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
install(TARGETS 
  controller
  commander
  terminal
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch urdf worlds config  DESTINATION share/${PROJECT_NAME})
ament_package()
