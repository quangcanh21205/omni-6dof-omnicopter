cmake_minimum_required(VERSION 3.8)
project(omni_offboard_cpp)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_msgs REQUIRED)

# Optional: Simulink-Coder-generated sources dropped into generated/
file(GLOB GEN_SRCS ${CMAKE_CURRENT_SOURCE_DIR}/generated/*.cpp)

add_executable(offboard_6dof_cpp
  src/offboard_6dof_cpp.cpp
  src/controller_glue.cpp
  ${GEN_SRCS})
target_include_directories(offboard_6dof_cpp PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/generated>)
ament_target_dependencies(offboard_6dof_cpp rclcpp px4_msgs)

# generated/ is populated (Simulink Coder output, self-contained incl. tmwtypes.h)
# and glue is wired -> use the generated controller instead of the fallback.
target_compile_definitions(offboard_6dof_cpp PRIVATE USE_SIMULINK_CODEGEN)

install(TARGETS offboard_6dof_cpp DESTINATION lib/${PROJECT_NAME})
ament_package()
