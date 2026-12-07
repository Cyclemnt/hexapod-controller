cmake_minimum_required(VERSION 3.16)
project(hexapod_hardware)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Werror)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/posix_serial_port.cpp
  src/sts3215_protocol.cpp
  src/sts3215_bus.cpp
  src/hexapod_system_hardware.cpp
  src/posix_i2c_bus.cpp
  src/bno055_driver.cpp
  src/bno055_imu_node.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  rclcpp_lifecycle
  sensor_msgs
  diagnostic_msgs
  realtime_tools
  hardware_interface
  pluginlib
)

add_executable(bno055_imu_node
  src/bno055_imu_main.cpp
)
target_link_libraries(bno055_imu_node ${PROJECT_NAME})
ament_target_dependencies(bno055_imu_node
  rclcpp
  sensor_msgs
)

pluginlib_export_plugin_description_file(hardware_interface hexapod_hardware.xml)

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS bno055_imu_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(FILES hexapod_hardware.xml
  DESTINATION share/${PROJECT_NAME}
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp rclcpp_lifecycle sensor_msgs diagnostic_msgs realtime_tools hardware_interface pluginlib)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  set(ament_cmake_uncrustify_FOUND TRUE)
  set(ament_cmake_flake8_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  ament_add_gtest(test_sts3215_protocol test/test_sts3215_protocol.cpp)
  target_link_libraries(test_sts3215_protocol ${PROJECT_NAME})

  ament_add_gtest(test_hexapod_hardware_interface test/test_hexapod_hardware_interface.cpp)
  target_link_libraries(test_hexapod_hardware_interface ${PROJECT_NAME})

  ament_add_gtest(test_bno055_driver test/test_bno055_driver.cpp)
  target_link_libraries(test_bno055_driver ${PROJECT_NAME})
endif()

ament_package()
