cmake_minimum_required(VERSION 3.8)
project(robot_patrol)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(get_direction_srv REQUIRED)

add_executable(patrol_with_service src/patrol_with_service.cpp)
ament_target_dependencies(patrol_with_service
  rclcpp
  get_direction_srv
  sensor_msgs
)

add_executable(direction_service src/direction_service.cpp)
ament_target_dependencies(direction_service
  rclcpp
  get_direction_srv
  std_msgs
  sensor_msgs
  geometry_msgs
)

add_executable(test_direction_service src/test_service.cpp)
ament_target_dependencies(test_direction_service
  rclcpp
  get_direction_srv
  std_msgs
  sensor_msgs)

#Create executables
add_executable(patrol src/patrol.cpp)
ament_target_dependencies(patrol rclcpp)

# Specify libraries to link a library or executable target against
ament_target_dependencies(patrol
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
  get_direction_srv
)



#Install executables
install(TARGETS  patrol direction_service test_direction_service patrol_with_service
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files
install(DIRECTORY
  launch
  rviz
  DESTINATION share/${PROJECT_NAME}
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
