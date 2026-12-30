cmake_minimum_required(VERSION 3.20)
project(hexapod_controller)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic -Werror)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(hexapod_core REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(locomotion_engine_node
    src/locomotion_engine_node.cpp
)
target_include_directories(locomotion_engine_node PRIVATE include)
ament_target_dependencies(locomotion_engine_node
    rclcpp
    geometry_msgs
    std_msgs
    sensor_msgs
    std_srvs
    hexapod_core
    nav_msgs
    tf2_ros
)

install(TARGETS locomotion_engine_node
    RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch
    DESTINATION share/${PROJECT_NAME}
)

ament_package()
