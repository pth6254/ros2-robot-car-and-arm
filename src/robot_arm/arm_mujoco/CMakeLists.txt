cmake_minimum_required(VERSION 3.8)
project(arm_mujoco)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS
  scripts/generate_mjcf.py
  scripts/record_response.py
  scripts/compare_responses.py
  scripts/identify_servo.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
