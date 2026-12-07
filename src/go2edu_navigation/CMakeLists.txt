cmake_minimum_required(VERSION 3.8)
project(go2edu_navigation)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY
    behavior_trees
    config
    launch
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/dynamic_obstacle_costmap_bridge.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_nav2_configs test/test_nav2_configs.py)
endif()

ament_package()
