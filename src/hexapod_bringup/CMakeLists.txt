cmake_minimum_required(VERSION 3.8)
project(hexapod_bringup)

# find dependencies
find_package(ament_cmake REQUIRED)

# Install launch files and config directories
install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.py" PATTERN "*.yaml"
)

# Install Python teleop executable
install(PROGRAMS
  scripts/teleop_keyboard.py
  scripts/contact_model.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME teleop_keyboard
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
