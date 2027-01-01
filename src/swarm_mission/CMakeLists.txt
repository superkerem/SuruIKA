cmake_minimum_required(VERSION 3.20)
project(swarm_mission NONE)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/mission_node scripts/demo_operator_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_state_machine test/test_state_machine.py)
  ament_add_pytest_test(test_station test/test_station.py)
endif()

ament_package()
