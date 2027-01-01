cmake_minimum_required(VERSION 3.20)
project(swarm_coordination NONE)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/coordination_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_election test/test_election.py)
  ament_add_pytest_test(test_formation test/test_formation.py)
endif()

ament_package()
