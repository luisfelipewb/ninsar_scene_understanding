cmake_minimum_required(VERSION 3.16)
project(ninsar_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config rviz DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_dynamic_classes test/test_dynamic_classes.py)
endif()

ament_package()
