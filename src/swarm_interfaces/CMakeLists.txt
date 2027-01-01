cmake_minimum_required(VERSION 3.20)
project(swarm_interfaces)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ElectionMessage.msg"
  "msg/GridCell.msg"
  "msg/Heartbeat.msg"
  "msg/LeaderAnnouncement.msg"
  "msg/MapUpdate.msg"
  "msg/MissionState.msg"
  "msg/MissionStatus.msg"
  "msg/MissionTarget.msg"
  "msg/SwarmEvent.msg"
  "srv/StartMission.srv"
  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs
)

install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_message_contract test/test_message_contract.py)
  ament_add_pytest_test(test_topic_contract test/test_topic_contract.py TIMEOUT 120)
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
