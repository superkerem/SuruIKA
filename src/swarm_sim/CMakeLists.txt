cmake_minimum_required(VERSION 3.20)
project(swarm_sim)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(webots_ros2_driver REQUIRED)

add_library(swarm_hal_core STATIC src/hal_core.cpp)
target_include_directories(swarm_hal_core PUBLIC include)
target_compile_options(swarm_hal_core PRIVATE -Wall -Wextra -Wpedantic)
set_target_properties(swarm_hal_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_library(swarm_sim_plugins SHARED src/swarm_robot_driver.cpp src/simulation_supervisor.cpp)
target_include_directories(swarm_sim_plugins PRIVATE include)
target_link_libraries(swarm_sim_plugins swarm_hal_core)
ament_target_dependencies(swarm_sim_plugins
  geometry_msgs
  nav_msgs
  pluginlib
  rclcpp
  rosgraph_msgs
  sensor_msgs
  std_msgs
  webots_ros2_driver
)
pluginlib_export_plugin_description_file(webots_ros2_driver swarm_sim_plugins.xml)

install(TARGETS swarm_sim_plugins
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY protos urdf DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/generate_scenario DESTINATION lib/${PROJECT_NAME})
ament_python_install_package(${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_gtest(test_hal_core test/test_hal_core.cpp)
  target_link_libraries(test_hal_core swarm_hal_core)
  ament_add_pytest_test(test_scenario test/test_scenario.py TIMEOUT 300)
  ament_add_pytest_test(test_robot_model test/test_robot_model.py)
endif()

ament_package()
