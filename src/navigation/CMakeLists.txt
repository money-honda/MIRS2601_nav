cmake_minimum_required(VERSION 3.8)
project(navigation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# 必要に応じて他の依存パッケージを追加
# find_package(nav2_amcl REQUIRED)
# find_package(nav2_map_server REQUIRED)
# find_package(nav2_planner REQUIRED)
# find_package(nav2_controller REQUIRED)
# find_package(nav2_lifecycle_manager REQUIRED)
# find_package(robot_state_publisher REQUIRED)
# find_package(joint_state_publisher_gui REQUIRED)
# find_package(tf2_ros REQUIRED)

# build テスト用
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

# install ディレクトリに launch, config, maps をコピーする
install(
  DIRECTORY launch config maps urdf rviz
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/fake_navigate_to_pose.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME fake_navigate_to_pose
)

install(
  PROGRAMS
    scripts/mirs_patrol.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME mirs_patrol
)

install(
  PROGRAMS
    scripts/virtual_mirs_robot.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME virtual_mirs_robot
)

install(
  PROGRAMS
    scripts/dummy_lidar.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME dummy_lidar
)

install(
  PROGRAMS
    scripts/scan_self_filter.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME scan_self_filter
)

# ament_package は必須
ament_package()
