cmake_minimum_required(VERSION 3.15)
project(smooth_calib_consumer)

find_package(smooth_calib CONFIG REQUIRED)
add_executable(consumer main.cpp)
target_link_libraries(consumer PRIVATE smooth::calib)
