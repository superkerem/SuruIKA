cmake_minimum_required(VERSION 3.20)
project(swarm_bringup NONE)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  ament_add_pytest_test(test_local_minimum_chain test/test_local_minimum_chain.py TIMEOUT 120)
  ament_add_pytest_test(test_node_startup test/test_node_startup.py TIMEOUT 120)
  add_launch_test(test/test_swarm_integration.py TIMEOUT 300)
  ament_add_pytest_test(test_parameters test/test_parameters.py)
endif()

ament_package()
