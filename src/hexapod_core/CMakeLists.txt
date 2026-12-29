cmake_minimum_required(VERSION 3.20)
project(hexapod_core)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic -Werror)
endif()

find_package(ament_cmake REQUIRED)

add_library(${PROJECT_NAME}
    src/kinematics/analytical_leg_kinematics.cpp
    src/actuator/joint.cpp
    src/robot/leg.cpp
    src/robot/hexapod_geometry.cpp
    src/locomotion/swing_trajectory_generator.cpp
    src/locomotion/gait_scheduler.cpp
    src/locomotion/contact_detector.cpp
    src/locomotion/leg_locomotion_controller.cpp
    src/locomotion/terrain_estimator.cpp
    src/locomotion/locomotion_engine.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})

install(DIRECTORY include/
    DESTINATION include/${PROJECT_NAME}
)

install(TARGETS ${PROJECT_NAME}
    EXPORT export_${PROJECT_NAME}
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
    INCLUDES DESTINATION include/${PROJECT_NAME}
)

ament_package()
