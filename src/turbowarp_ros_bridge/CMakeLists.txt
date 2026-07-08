cmake_minimum_required(VERSION 3.8)
project(turbowarp_ros_bridge)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(
  FILES WEBSOCKET_PROTOCOL.md
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/ws_gateway.py
    scripts/send_test_message.py
    scripts/turbowarp_command_node.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
