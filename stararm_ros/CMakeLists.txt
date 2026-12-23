cmake_minimum_required(VERSION 3.22)
project(stararm_ros)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_tools_node test/test_tools_node.py TIMEOUT 180)
  ament_add_pytest_test(test_follower_sim test/test_follower_sim.py TIMEOUT 90)
  ament_add_pytest_test(test_leader_reader test/test_leader_reader.py TIMEOUT 60)
endif()

ament_package()
