cmake_minimum_required(VERSION 3.8)
project(reactive_nav)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/SensorFrame.msg"
  DEPENDENCIES std_msgs
)

add_executable(controller_node
  src/controller_node.cpp
  apf/apf_core.c
  apf/apf_controller.c)
target_include_directories(controller_node PRIVATE apf include)
ament_target_dependencies(controller_node
  rclcpp
  geometry_msgs
  std_msgs)

rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(controller_node "${cpp_typesupport_target}")

install(TARGETS controller_node
  DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS scripts/sensor_packer_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME sensor_packer_node)

install(PROGRAMS scripts/stm32_cmd_vel_watchdog.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME stm32_cmd_vel_watchdog)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/)
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}/)

ament_export_dependencies(rosidl_default_runtime std_msgs)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
