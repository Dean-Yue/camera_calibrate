cmake_minimum_required(VERSION 3.10)
project(camera_calibrate)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(OpenCV REQUIRED)

include_directories(
    ${OpenCV_INCLUDE_DIRS}
    ${CMAKE_CURRENT_SOURCE_DIR}
)

add_executable(camera_calibrate_node
    camera_calibrate_node.cpp
    camera_calibrate.cpp
)

target_link_libraries(camera_calibrate_node
    ${OpenCV_LIBS}
)
