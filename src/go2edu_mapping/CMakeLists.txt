cmake_minimum_required(VERSION 3.8)
project(go2edu_mapping)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY
    config
    launch
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/map_quality_evaluator.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_map_quality_evaluator test/test_map_quality_evaluator.py)
endif()

ament_package()
