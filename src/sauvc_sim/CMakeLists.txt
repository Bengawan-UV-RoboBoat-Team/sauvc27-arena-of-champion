cmake_minimum_required(VERSION 3.16)
project(sauvc_sim)

find_package(ament_cmake REQUIRED)

# tools: launch memakai floor_z() dari tools/generate_pool.py
install(DIRECTORY launch config worlds models tools
  DESTINATION share/${PROJECT_NAME})

# source install/setup.bash -> model://... di models/ bisa ditemukan Gazebo
# Node Python: pembiasan kamera bawah air & perekam kamera
install(PROGRAMS nodes/underwater_camera.py nodes/camera_recorder.py DESTINATION lib/${PROJECT_NAME})

ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/${PROJECT_NAME}.dsv.in")

ament_package()
