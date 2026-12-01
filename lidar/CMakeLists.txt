cmake_minimum_required(VERSION 3.16)
project(robot_lidar_tcp)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/bin)
# --- Unitree SDK ---
include_directories(${CMAKE_SOURCE_DIR}/unitree_lidar_sdk/include)
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/core)
link_directories(${CMAKE_SOURCE_DIR}/unitree_lidar_sdk/lib/${CMAKE_SYSTEM_PROCESSOR})

# Zone 1: Pure LiDAR acquisition + raw SHM writer + L2RAW01 + deterministic DISTANCE watchdog (port 9002)
add_executable(robot_lidar_tcp robot_lidar_tcp.cpp)
target_link_libraries(robot_lidar_tcp PRIVATE pthread unilidar_sdk2 zmq rt)
target_include_directories(robot_lidar_tcp PRIVATE /usr/include/eigen3 ${CMAKE_CURRENT_SOURCE_DIR}/core)

# Zone 2a: Isolated LIDAR-PROC service (deskewing + SurfacePatch + LIDAR-ODO, port 9224)
add_executable(lidar_proc_service lidar_proc_service.cpp)
target_include_directories(lidar_proc_service PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/core)
target_link_libraries(lidar_proc_service PRIVATE pthread zmq rt)
target_compile_options(lidar_proc_service PRIVATE -O3 -Wall -Wextra)

add_executable(lidar_replay tools/lidar_replay.cpp)
target_include_directories(lidar_replay PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/core)
target_compile_options(lidar_replay PRIVATE -O3 -Wall -Wextra)

add_executable(test_lidar_core tools/test_lidar_core.cpp)
target_include_directories(test_lidar_core PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/core)
target_compile_options(test_lidar_core PRIVATE -O3 -Wall -Wextra)
