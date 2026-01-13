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
