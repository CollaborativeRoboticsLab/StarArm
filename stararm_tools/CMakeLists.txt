cmake_minimum_required(VERSION 3.8)
project(stararm_tools)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(stararm_msgs REQUIRED)

add_executable(stararm_tools_node src/stararm_tools.cpp)
target_compile_features(stararm_tools_node PUBLIC c_std_99 cxx_std_17)
ament_target_dependencies(
  stararm_tools_node
  "moveit_ros_planning_interface"
  "rclcpp"
  "rcl_interfaces"
  "geometry_msgs"
  "sensor_msgs"
  "stararm_msgs"
)
add_executable(topic_publisher src/topic_publisher.cpp)
target_compile_features(topic_publisher PUBLIC c_std_99 cxx_std_17)
ament_target_dependencies(topic_publisher rclcpp geometry_msgs stararm_msgs)

install(TARGETS stararm_tools_node topic_publisher
  DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/leader_follower_preview.py scripts/leader_joint_state_relay.py
  DESTINATION lib/${PROJECT_NAME})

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
