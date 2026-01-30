cmake_minimum_required(VERSION 3.8)
project(qp_ik_solver)

set(CMAKE_CXX_STANDARD 17)

# ------------------------
# Dependencies
# ------------------------
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OsqpEigen REQUIRED)
find_package(osqp REQUIRED)

# ------------------------
# IK library
# ------------------------
add_library(${PROJECT_NAME}_lib
  src/ik_solver.cpp
  src/qp_ik_solver.cpp
)
# Make sure the library is position-independent (required when linking
# a static archive into a shared object such as a Python extension)
set_target_properties(${PROJECT_NAME}_lib PROPERTIES POSITION_INDEPENDENT_CODE ON)

target_include_directories(${PROJECT_NAME}_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${PROJECT_NAME}_lib
  rclcpp
  orocos_kdl
  kdl_parser
  Eigen3
  OsqpEigen
)

target_link_libraries(${PROJECT_NAME}_lib
  OsqpEigen::OsqpEigen
  osqp
  ${KDL_LIBRARIES}
)

# ------------------------
# Demo executable
# ------------------------
add_executable(ik_demo examples/test_qp_ik.cpp)
target_link_libraries(ik_demo ${PROJECT_NAME}_lib OsqpEigen::OsqpEigen osqp)
ament_target_dependencies(ik_demo
  rclcpp
  orocos_kdl
  kdl_parser
  Eigen3
)

# ------------------------
# Python bindings (pybind11)
# ------------------------
# Ensure a Python dev environment is found before asking pybind11 to create modules
find_package(Python3 REQUIRED COMPONENTS Interpreter Development)
find_package(pybind11 REQUIRED)
pybind11_add_module(qp_kdl_ik python_bindings/pybind_ik.cpp)

target_include_directories(qp_kdl_ik PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_link_libraries(qp_kdl_ik PRIVATE ${PROJECT_NAME}_lib)
# Note: avoid calling ament_target_dependencies here because it uses the plain
# form of target_link_libraries while pybind11/FindPython already used the
# keyword form; mixing them causes a CMake error. The needed deps are
# transitively linked via ${PROJECT_NAME}_lib.

# Install python module
install(TARGETS qp_kdl_ik
  LIBRARY DESTINATION lib
)

# ------------------------
# Install
# ------------------------
install(TARGETS ${PROJECT_NAME}_lib ik_demo
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}   # ✅ 可执行文件放这里
)

install(DIRECTORY include/ DESTINATION include)

# ------------------------
# Export for ROS2
# ------------------------
ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME}_lib)
ament_export_dependencies(rclcpp orocos_kdl kdl_parser Eigen3 OsqpEigen osqp)

ament_package()
