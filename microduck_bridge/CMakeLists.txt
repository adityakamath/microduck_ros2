cmake_minimum_required(VERSION 3.28)
project(microduck_bridge)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/AudioFrame.msg"
  "msg/JointTelemetry.msg"
  DEPENDENCIES std_msgs
)
ament_python_install_package(microduck_bridge_node)
# Preserve the ROS and media library paths through launch on macOS, where /usr/bin/env strips them.
configure_file(scripts/microduck_bridge.in microduck_bridge @ONLY)
install(PROGRAMS "${CMAKE_CURRENT_BINARY_DIR}/microduck_bridge" DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
ament_export_dependencies(rosidl_default_runtime)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_bridge test
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
  )
endif()

ament_package()
