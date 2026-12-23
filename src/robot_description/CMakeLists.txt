cmake_minimum_required(VERSION 3.8)
project(robot_description)

find_package(ament_cmake REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

set(gemini_mesh "${CMAKE_CURRENT_BINARY_DIR}/gemini_335l.dae")
add_custom_command(
  OUTPUT "${gemini_mesh}"
  COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/scripts/gemini_335l.py" "${gemini_mesh}"
  DEPENDS scripts/gemini_335l.py
  VERBATIM
)
add_custom_target(gemini_visual ALL DEPENDS "${gemini_mesh}")
install(FILES "${gemini_mesh}" DESTINATION share/${PROJECT_NAME}/meshes)

install(
  DIRECTORY urdf
  DESTINATION share/${PROJECT_NAME}
)

install(
  FILES README.md
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
