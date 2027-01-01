cmake_minimum_required(VERSION 3.20)
project(swarm_ground_station)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(std_srvs REQUIRED)
find_package(swarm_interfaces REQUIRED)

if(TARGET Qt6::Widgets)
  set(QT_WIDGETS Qt6::Widgets)
else()
  find_package(Qt5 REQUIRED COMPONENTS Widgets)
  set(QT_WIDGETS Qt5::Widgets)
endif()

add_library(swarm_mission_panel SHARED
  include/swarm_ground_station/mission_panel.hpp
  src/mission_panel.cpp
)
set_target_properties(swarm_mission_panel PROPERTIES AUTOMOC ON)
target_include_directories(swarm_mission_panel PRIVATE include)
target_compile_definitions(swarm_mission_panel PRIVATE QT_NO_KEYWORDS)
ament_target_dependencies(swarm_mission_panel
  geometry_msgs
  pluginlib
  rclcpp
  rviz_common
  std_srvs
  swarm_interfaces
)
target_link_libraries(swarm_mission_panel ${QT_WIDGETS})
pluginlib_export_plugin_description_file(rviz_common swarm_ground_station_plugins.xml)

install(TARGETS swarm_mission_panel
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY rviz DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/ground_station_node scripts/display_node DESTINATION lib/${PROJECT_NAME})
ament_python_install_package(${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_mission_desk test/test_mission_desk.py)
  ament_add_pytest_test(test_scene test/test_scene.py)
endif()

ament_package()
