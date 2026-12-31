cmake_minimum_required(VERSION 3.16)
project(xiaolan_yolo_detection)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/PerceptionStatus.msg" "msg/XiaolanDetection.msg"
  "msg/XiaolanTarget.msg" "msg/TagDetection.msg"
  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs)
ament_export_dependencies(rosidl_default_runtime)

# rosidl owns the xiaolan_yolo_detection Python namespace.
ament_get_python_install_dir(python_dir)
install(DIRECTORY xiaolan_ros DESTINATION "${python_dir}" PATTERN "__pycache__" EXCLUDE)
install(FILES models/best.onnx DESTINATION share/${PROJECT_NAME}/models)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/build_detector_engine scripts/record_tag_reference scripts/xiaolan_yolo_node scripts/xiaolan_target_3d_node scripts/xiaolan_tag_node
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  ament_add_pytest_test(test_tag_reference test/test_tag_reference.py TIMEOUT 45)
  ament_add_pytest_test(native test/test_native.py)
  ament_add_pytest_test(vision test/test_vision.py)
  add_launch_test(test/test_localization.py TIMEOUT 60)
endif()
ament_package()
