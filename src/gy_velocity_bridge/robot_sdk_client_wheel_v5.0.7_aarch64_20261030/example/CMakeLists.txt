cmake_minimum_required(VERSION 3.16)
project(robot_sdk_demo_customer LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)

set(SDK_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/..")

add_executable(robot_sdk_demo robot_sdk_demo.cpp)
target_include_directories(robot_sdk_demo PRIVATE "${SDK_ROOT}/include")
target_link_libraries(robot_sdk_demo PRIVATE
  "${SDK_ROOT}/lib/libCrobotcontroller.so"
  Threads::Threads)
find_package(Threads REQUIRED)

# 运行时: export LD_LIBRARY_PATH=../lib:$LD_LIBRARY_PATH
# 局域网: export FASTRTPS_DEFAULT_PROFILES_FILE=../config/fastdds_no_shm.xml
