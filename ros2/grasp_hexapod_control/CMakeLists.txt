cmake_minimum_required(VERSION 3.16)
project(grasp_hexapod_control)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d imgcodecs)
find_package(yaml-cpp REQUIRED)
find_package(grasp_hexapod_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_library(grasp_hexapod_control_core STATIC
  src/math_utils.cpp
  src/kinematics.cpp
  src/config_io.cpp
  src/climb_compact.cpp
  src/approach_mode.cpp
  src/climb_mode.cpp
  src/dock_mode.cpp
  src/control.cpp
)
target_compile_features(grasp_hexapod_control_core PUBLIC cxx_std_17)
target_include_directories(grasp_hexapod_control_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/vendor>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(grasp_hexapod_control_core PUBLIC Eigen3::Eigen yaml-cpp)

# Preserve the bit-exact FK regression on Jetson. GCC contraction and Eigen 3.4's
# explicit NEON FMA intrinsic both change rounding. Inline Eigen callers need
# the same options as the core.
if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$"
    AND CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
  target_compile_options(grasp_hexapod_control_core PUBLIC -ffp-contract=off -U__ARM_FEATURE_FMA)
endif()

add_library(grasp_hexapod_ring_core STATIC
  src/ring_detection.cpp
  src/ring_dock_mode.cpp)
target_compile_options(grasp_hexapod_ring_core PRIVATE -ffp-contract=off)
target_link_libraries(grasp_hexapod_ring_core PUBLIC grasp_hexapod_control_core ${OpenCV_LIBS})
set_target_properties(grasp_hexapod_control_core grasp_hexapod_ring_core
  PROPERTIES POSITION_INDEPENDENT_CODE ON)
install(TARGETS grasp_hexapod_control_core grasp_hexapod_ring_core
  EXPORT export_${PROJECT_NAME} ARCHIVE DESTINATION lib)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 yaml-cpp OpenCV)

install(DIRECTORY include/grasp_hexapod_control_cpp vendor/nlohmann DESTINATION include/${PROJECT_NAME})

add_executable(preview_node src/preview_node.cpp)
ament_target_dependencies(preview_node ament_index_cpp grasp_hexapod_msgs rcl_interfaces rclcpp sensor_msgs)
target_link_libraries(preview_node grasp_hexapod_control_core)
install(TARGETS preview_node DESTINATION lib/${PROJECT_NAME})
install(FILES test/ring_fixtures/full.png DESTINATION share/${PROJECT_NAME}/fixtures)
install(DIRECTORY launch rviz DESTINATION share/${PROJECT_NAME})
install(FILES
  config/climb_compact.json
  config/climb_front_v16_7.json
  config/dock_camera.yaml
  config/dock_system.yaml
  config/workspace_bounds.csv
  DESTINATION share/${PROJECT_NAME}/config)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  foreach(test IN ITEMS
      test_kinematics_golden test_walk_guard test_knee_sag_comp
      test_climb_joint_space test_golden_config test_golden_trajectory)
    ament_add_gtest(${test} test/${test}.cpp)
    target_link_libraries(${test} grasp_hexapod_control_core)
    target_compile_definitions(${test} PRIVATE
      GRASP_CONTROL_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config"
      GRASP_GOLDEN_JSON="${CMAKE_CURRENT_SOURCE_DIR}/test/golden_control_trajectories.json")
  endforeach()
  find_package(grasp_hexapod_description REQUIRED)
  get_filename_component(description_share "${grasp_hexapod_description_DIR}" DIRECTORY)
  target_compile_definitions(test_golden_config PRIVATE
    GRASP_DESCRIPTION_MESH_DIR="${description_share}/meshes")
  ament_add_gtest(test_ring_native test/test_ring_native.cpp)
  target_link_libraries(test_ring_native grasp_hexapod_ring_core)
  target_compile_definitions(test_ring_native PRIVATE
    RING_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config"
    RING_FIXTURE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/ring_fixtures"
    RING_FIXTURE_JSON="${CMAKE_CURRENT_SOURCE_DIR}/test/ring_fixtures/expected.json")

  add_launch_test(test/test_preview.py TARGET preview_stand TIMEOUT 45)
  add_launch_test(test/test_preview.py TARGET preview_walk TIMEOUT 45 ARGS demo_walk:=true)
  set_tests_properties(preview_stand preview_walk PROPERTIES RUN_SERIAL TRUE)
endif()

ament_package()
