cmake_minimum_required(VERSION 3.16)
project(grasp_hexapod_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/SensorHealth.msg"
  "msg/SensorHealthArray.msg"
  "msg/RemoteCmd.msg"
  "msg/EncoderState.msg"
  "msg/BtNodeState.msg"
  "msg/BtStateArray.msg"
  "msg/ModeStatus.msg"
  "srv/SwitchMode.srv"
  "srv/GripperAct.srv"
  "srv/SimInject.srv"
  DEPENDENCIES std_msgs
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(interfaces test/test_interfaces.py)
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
