cmake_minimum_required(VERSION 3.16)
project(sauvc_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config worlds models
  DESTINATION share/${PROJECT_NAME})

# source install/setup.bash -> model://... di models/ bisa ditemukan Gazebo
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/${PROJECT_NAME}.dsv.in")

ament_package()
