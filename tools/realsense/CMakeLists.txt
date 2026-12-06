cmake_minimum_required(VERSION 3.16)
project(realsense_communication_tests LANGUAGES CXX)

find_package(realsense2 CONFIG REQUIRED)

foreach(program rs_receive rs_send)
    add_executable(${program} ${program}.cpp)
    target_compile_features(${program} PRIVATE cxx_std_17)
    target_link_libraries(${program} PRIVATE realsense2::realsense2)
    target_compile_options(${program} PRIVATE -Wall -Wextra -Wpedantic)
endforeach()
