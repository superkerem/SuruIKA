cmake_minimum_required(VERSION 3.20)
project(swarm_common NONE)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_common test/test_common.py)
  ament_add_pytest_test(test_ros_contract test/test_ros_contract.py)
endif()

ament_package()
